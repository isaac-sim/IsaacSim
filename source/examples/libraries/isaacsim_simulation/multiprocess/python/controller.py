# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""The controller's process: step the 30 Hz controller the host attached, through the host's simulation server."""

from __future__ import annotations

import argparse
import contextlib

from isaacsim.common.exceptions import StatusError
from isaacsim.context.remote import RemoteExecutionEndpoint, RemoteExecutionEndpointConfig
from isaacsim.simulation import SimulationView
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig

# The identifier the host serves its simulation under, as in main.py.
SIMULATION_ID = "multiprocess"


def main() -> None:
    """Step the controller from its own process."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("address", metavar="HOST:PORT", help="Address of the host's simulation server.")
    address = parser.parse_args().address
    # The endpoint calls the host over a gRPC connection, and names the simulation and the participant the host
    # attached; the host decides its rate.
    connection = GrpcConnection.create(GrpcConnectionConfig(address))
    endpoint = RemoteExecutionEndpoint.connect(RemoteExecutionEndpointConfig(connection, SIMULATION_ID, "controller"))
    # The same SimulationView an in-process component uses, so the loop below is unchanged.
    controller = SimulationView.create(endpoint)
    activations = 0
    try:
        while controller.step():
            command = int(controller.read("/Sensor", "observation").numpy()[0]) * 10
            controller.write("/Controller", "command", [command])
            print(f"{controller.current_time} ns controller: command={command}", flush=True)
            activations += 1
    except Exception as error:
        # Tell the host, so the run fails now instead of waiting for this participant. The run may already have
        # ended, so a failed report keeps the original error.
        with contextlib.suppress(StatusError):
            endpoint.participant_failed(str(error))
        raise
    print(f"controller={activations} activations", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
