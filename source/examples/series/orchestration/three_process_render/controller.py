# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""The controller's process: run the host's simulation for one second, then stop it."""

from __future__ import annotations

import argparse
import os

from isaacsim.context.remote import make_remote_context
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig
from scene import DURATION_NS, SIMULATION_ID, TOKEN_VARIABLE


def main() -> None:
    """Step the host's run and stop it, from a process without a stage or participants.

    Raises:
        StatusError: The host refused a command or the run failed.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("address", metavar="HOST:PORT", help="Address of the host's simulation server.")
    address = parser.parse_args().address
    # Without a stage the context only joins the simulation, whose run commands go to the host.
    connection = GrpcConnection.create(GrpcConnectionConfig(address))
    simulation = make_remote_context(connection, SIMULATION_ID, access_token=os.environ[TOKEN_VARIABLE]).simulation
    simulation.create()
    try:
        # Playing right away is safe: the host's time zero waits for the renderer to join and initialize.
        simulation.step(DURATION_NS)
        print(f"Controller ran the simulation to {simulation.current_time} ns.", flush=True)
    finally:
        # Stop ends the host's run normally: the renderer sees it end and finishes, and so does the host.
        simulation.stop()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
