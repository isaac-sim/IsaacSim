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

"""Simulate one contact sensor on a falling cube with ovsensors, run as a simulation participant.

The sensor is an ``IsaacContactSensor`` prim authored through the client API as a child of the rigid cube that it reads.
The cube falls onto a ground plane. The simulation runs a physics participant and a sensor participant, in that order,
and ``main()`` prints the latest sample every quarter second.

``--engine`` selects the physics engine, ``physx`` (the default) or ``newton``. The sensor is the same for both.
"""

from __future__ import annotations

import argparse
import gc
from contextlib import ExitStack

# Import Isaac Sim's native libraries first. They need Isaac Sim's OpenUSD build loaded before any other, including
# `pxr` and the physics engines.
import isaacsim.usd.ovstage  # noqa: F401
import numpy as np
from isaacsim.client.prims import Prim
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.physics_scenes import PhysicsScene
from isaacsim.client.prims.sensors.physics import ContactSensor
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.physics.manager import PhysicsConfig, PhysicsManager, make_physics
from isaacsim.sensors.outputs import OutputSelection, read_output_frames
from isaacsim.sensors.participant import make_participant
from isaacsim.sensors.physics.sensor import PROVIDER_TOKEN, Contact, make_physics_provider
from isaacsim.simulation import IParticipant, RationalRate, make_simulation

ENGINES = ("physx", "newton")
DEFAULT_ENGINE = "physx"

# The sensor is a child of the cube that it reads. The cube starts one meter above the ground, so it lands about 0.45
# seconds into the run, and then rests on the ground.
CUBE = "/World/Cube"
SENSOR_PATH = f"{CUBE}/ContactSensor"
CUBE_SIZE = 1.0
CUBE_MASS = 1.0  # kg
DROP_HEIGHT = CUBE_SIZE / 2 + 1.0  # m

# Physics and the sensor participant run at 60 Hz. The participant sits right after physics (positions 1 and 2), so it
# reads the engine's latest contacts, and the impulse of a contact is its force times that step. The sensor itself can
# sample at a lower rate than the participant.
RATE_HZ = 60
REPORT_INTERVAL_NS = 250_000_000
REPORTS = 8

# The sensor reports the force magnitude and whether the cube is in contact, and the contacts themselves: their
# position and the impulse that each applies to the cube in one step.
OUTPUT_NAMES = (ContactSensor.FORCE_MAGNITUDE, ContactSensor.IN_CONTACT, ContactSensor.CONTACTS)
CONTACT_CHANNELS = (ContactSensor.POSITION_CHANNEL, ContactSensor.IMPULSE_CHANNEL)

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
        from isaacsim.physics_engines.newton import MuJoCoSolverConfig, NewtonConfig

        config.engine_config = NewtonConfig(device="cpu", solver=MuJoCoSolverConfig())
    physics = make_physics(config)
    if not PhysicsManager.get_instance().switch_physics_engine(engine):
        physics.close()
        raise RuntimeError(f"The {engine} physics engine is unavailable.")
    return physics


def _author_scene(stage: LocalContext, sensor_rate_hz: float) -> list[str]:
    """Author a ground plane, a rigid cube and a contact sensor on the cube, and return the sensor's product path.

    Args:
        stage: The local context, before it is finalized.
        sensor_rate_hz: Rate at which the sensor samples.

    Returns:
        The RenderProduct path of the sensor, in a list of one.
    """
    Stage(stage).define_prim("/World")
    GroundPlane.define(stage, "/World/Ground", sizes=100.0)
    Cube.define(stage, [CUBE], sizes=CUBE_SIZE).set_local_poses(translations=[[0.0, 0.0, DROP_HEIGHT]])
    PhysicsScene.define(stage, "/World/PhysicsScene")
    ColliderBody.apply(stage, [CUBE])
    body = RigidBody.apply(stage, [CUBE], masses=[[CUBE_MASS]])
    # A body that comes to rest falls asleep, and PhysX then reports no contacts for it. A sleep threshold of 0 keeps the
    # cube awake, so the sensor keeps reporting the cube's weight while it rests on the ground.
    body.set_sleep_thresholds(np.array([[0.0]]))
    # PhysX reports the contacts of the bodies that carry this schema. Newton reports them for any rigid body.
    Prim(stage, [CUBE]).apply_api("PhysxContactReportAPI")

    # Creates the sensor prim, a RenderProduct on it, and a RenderVar for each output.
    sensor = ContactSensor.define(
        stage,
        [SENSOR_PATH],
        outputs=list(OUTPUT_NAMES),
        output_channels={ContactSensor.CONTACTS: list(CONTACT_CHANNELS)},
        frame_rate=RationalRate.from_hz(sensor_rate_hz),
    )
    return sensor.get_render_products().paths


def _print_sample(context: LocalContext, product: str) -> bool:
    """Print the latest sample of the sensor: the force, whether the cube is in contact, and each contact.

    Args:
        context: The local context over the simulation's stage, read while the simulation is paused.
        product: The sensor's RenderProduct path.

    Returns:
        True if the sample was valid.
    """
    # One read takes the RenderVars' frames while nothing runs between steps, so they belong to the same step.
    frames = read_output_frames(context, [OutputSelection(f"{product}/{source}") for source in OUTPUT_NAMES]).frames
    if not all(frame.valid for frame in frames):
        print("t=  n/a    invalid  the sensor has no valid sample")
        return False
    force, in_contact, contacts = (frame.field().numpy() for frame in frames)
    # Contacts is shaped (N, C, 3): one row for each contact, and a vector of three for each of CONTACT_CHANNELS.
    contacts = contacts.reshape(-1, len(CONTACT_CHANNELS), 3)
    print(
        f"t={frames[0].end_time / 1e9:5.3f} s  in contact {bool(in_contact.reshape(-1)[0])!s:<5}"
        f"  force {force.reshape(-1)[0]:8.3f} N  contacts {len(contacts)}"
    )
    for position, impulse in contacts:
        print(f"    at {np.round(position, 3)}  impulse {np.round(impulse, 4)} N*s")
    return True


def main(engine: str = DEFAULT_ENGINE, sensor_rate_hz: float = RATE_HZ) -> None:
    """Run the example on ``engine``: drop the cube and print the samples of its contact sensor.

    Args:
        engine: The physics engine, ``"physx"`` or ``"newton"``.
        sensor_rate_hz: Rate at which the sensor samples, at most the 60 Hz of physics.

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
        products = _author_scene(stage, sensor_rate_hz)
        stage.finalize()

        valid_samples = 0
        simulation = None
        try:
            simulation = make_simulation(
                stage.stage_id, startup_timeout_ns=TIMEOUT_NS, activation_timeout_ns=TIMEOUT_NS
            )
            with simulation:
                simulation.create()

                # Attach the participants, physics first. Each runs on its own thread, paced by the
                # orchestrator. The sensor participant serves the contact sensor, and reads the cube's contacts
                # through `stage`.
                sensors = make_participant(
                    context=stage,
                    rate=RationalRate(RATE_HZ, 1),
                    name="isaacsim.example.contact",
                    # The participant serves the enabled RenderProducts whose provider token names its provider.
                    providers={PROVIDER_TOKEN: make_physics_provider(models=[Contact()])},
                )
                simulation.attach_participant("physics", physics, position=1)
                simulation.attach_participant("ovsensors", sensors, position=2)

                # Advance simulation time and read the sensor. Each `step()` blocks until the interval has
                # passed; the read then sees the latest value every participant wrote.
                try:
                    for _ in range(REPORTS):
                        simulation.step(REPORT_INTERVAL_NS)
                        valid_samples += _print_sample(stage, products[0])
                finally:
                    simulation.stop()
        finally:
            # Release the simulation, which borrows `stage`, before `stage` closes, also when the run failed.
            simulation = None

    print(f"Read {valid_samples} valid contact samples.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--engine", choices=ENGINES, default=DEFAULT_ENGINE, help="physics engine (default: physx)")
    parser.add_argument(
        "--sensor-rate", type=float, default=RATE_HZ, help=f"sensor sampling rate in Hz (default: {RATE_HZ})"
    )
    arguments = parser.parse_args()
    try:
        main(arguments.engine, arguments.sensor_rate)
    except KeyboardInterrupt:
        raise SystemExit(130) from None
