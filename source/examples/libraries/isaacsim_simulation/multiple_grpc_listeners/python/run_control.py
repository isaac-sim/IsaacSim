# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""The run-control process: step the host's run to 100 ms and stop it, through the host's control listener."""

from __future__ import annotations

import argparse

from isaacsim.context.remote import make_remote_context
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig

# The identifier the host serves its simulation under, as in main.py.
SIMULATION_ID = "multi_transport"


def main() -> None:
    """Join the host's simulation without a stage, step its run, and stop it."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("address", metavar="HOST:PORT", help="Address of the host's control listener.")
    address = parser.parse_args().address
    # Without a stage or participants, the context only joins the simulation, whose run commands go to the host.
    simulation = make_remote_context(GrpcConnection.create(GrpcConnectionConfig(address)), SIMULATION_ID).simulation
    simulation.create()
    # The run waits at each of the controller's activations for the controller, which steps through the other
    # listener, so this returns once the controller has stepped up to 100 ms.
    simulation.step_to(100_000_000)
    print(f"run control: stepped to {simulation.current_time} ns", flush=True)
    simulation.stop()
    simulation.wait()
    print("run control: stopped the run", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
