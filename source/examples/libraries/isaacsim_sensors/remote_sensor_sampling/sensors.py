# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""The sensor process: join the host's simulation and run the cube's IMU and contact sensor in it."""

from __future__ import annotations

import argparse
from contextlib import closing

# The sensor process imports Isaac Sim's native libraries first. They need Isaac Sim's OpenUSD build loaded before
# any other.
import isaacsim.usd.ovstage  # noqa: F401
from isaacsim.common.interfaces import IStage
from isaacsim.context.remote import make_remote_context
from isaacsim.sensors.participant import make_participant
from isaacsim.sensors.physics.sensor import PROVIDER_TOKEN, Contact, Imu, make_physics_provider
from isaacsim.simulation import IParticipant
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig
from scene import RATE, SENSOR_RATES_HZ, SIMULATION_ID, author_scene


def make_sensors(context: IStage) -> IParticipant:
    """Make the participant that runs both sensors, reading the cube through ``context``.

    The host calls this with its own ``LocalContext`` for ``--in-process``; the sensor process calls it with its
    ``RemoteContext``. Nothing else about the sensors differs.

    Args:
        context: The context the sensors read the cube's engine data through.

    Returns:
        A sensor participant at 60 Hz, to attach right after physics.
    """
    return make_participant(
        context=context,
        rate=RATE,
        name="remote_sensor_sampling.sensors",
        providers={PROVIDER_TOKEN: make_physics_provider(models=[Imu(), Contact()])},
    )


def main() -> None:
    """Author the host's scene, join its simulation, and run the sensors in the host's slot until the run ends.

    Raises:
        StatusError: The host refused to join this process or the run failed.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("address", metavar="HOST:PORT", help="Address of the host's simulation server.")
    parser.add_argument("--sensor-rate", type=int, choices=SENSOR_RATES_HZ, required=True, help="Sensor rate in Hz.")
    arguments = parser.parse_args()

    connection = GrpcConnection.create(GrpcConnectionConfig(arguments.address))
    context = make_remote_context(connection, SIMULATION_ID)
    context.create()
    with closing(context):
        # The sensors find their prims, products and parent body on this process's stage, so it holds the same scene.
        # Every value they sample is the host's: after finalize() the context reads it from the host.
        author_scene(context, arguments.sensor_rate)
        context.finalize()
        simulation = context.simulation
        simulation.create()
        # Attached as the host attached its slot: at 60 Hz, right after physics. Each read of the sensors is a plain
        # call of this context, which the host answers from its running engine while this slot runs.
        simulation.attach_participant("sensors", make_sensors(context), position=2)
        simulation.wait()
    print("Sensor process finished.", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
