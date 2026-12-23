# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""The sensor process of ``--placement remote``: join the benchmark's run and run its sensor participant there."""

from __future__ import annotations

import argparse
import json
import os
from contextlib import closing
from pathlib import Path

# Select the instrumentation before any import, as the benchmark does: durations for the phase report, and NVTX ranges
# for an Nsight trace.
import ovperf_collector as ovpc

ovpc.configure(modes=ovpc.InstrumentationMode.NVTX | ovpc.InstrumentationMode.RECORD)


def main() -> None:
    """Author the benchmark's scene, join its simulation, and run the sensor in its slot until the run ends.

    Raises:
        RuntimeError: The collector could not start.
    """
    # Imported after the collector is configured.
    from isaacsim.context.remote import make_remote_context
    from isaacsim.simulation import RationalRate
    from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig
    from workload import DEVICES, ENGINES, SENSORS, SIMULATION_ID, TIMEOUT_NS, author_scene, clock_offset, make_sensors

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("address", metavar="HOST:PORT", help="address of the benchmark's simulation server")
    parser.add_argument("--sensor", choices=SENSORS, required=True)
    parser.add_argument("--engine", choices=ENGINES, required=True)
    parser.add_argument("--physics-device", choices=DEVICES, required=True)
    parser.add_argument("--time-step", type=float, required=True)
    parser.add_argument("--sensor-rate", type=float, required=True)
    parser.add_argument("--capture", type=Path, help="save the recorded regions here, in seconds of the shared clock")
    args = parser.parse_args()

    # Native regions emit their NVTX ranges only in a process whose collector is initialized, as the benchmark's
    # always is; they record durations only while it collects.
    initialized = ovpc.init(component="benchmarks.sensors.physics.remote", gpu=False) == 0
    if args.capture is not None and (not initialized or ovpc.start_collection() != 0):
        raise RuntimeError(f"the collector did not start: {ovpc.get_last_error()}")
    # The same rates as the benchmark computes from the same options.
    rate = RationalRate.from_hz(1.0 / args.time_step)
    sensor_rate = RationalRate.from_hz(args.sensor_rate) if args.sensor_rate else rate
    context = make_remote_context(GrpcConnection.create(GrpcConnectionConfig(args.address)), SIMULATION_ID)
    context.create()
    with closing(context):
        # The sensor finds its prims and product on this process's stage; every value it samples is the benchmark's.
        author_scene(context, args.sensor, args.engine, args.physics_device, sensor_rate)
        context.finalize()
        simulation = context.simulation
        simulation.create()
        # A joined process does not learn the benchmark's activation limit, so the first frame is given three quarters
        # of it, as in the benchmark's process.
        sensors = make_sensors(context, args.sensor, rate, first_step_deadline=TIMEOUT_NS * 0.75e-9)
        simulation.attach_participant("ovsensors", sensors, position=2)
        simulation.wait()
    if args.capture is not None:
        offset = clock_offset()
        series = [entry for entry in ovpc.run()["series"] if entry["name"].startswith("scope.")]
        for entry in series:
            entry["t"] = [t + offset for t in entry["t"]]
        capture = {"pid": os.getpid(), "clock": "shared", "series": series}
        args.capture.write_text(json.dumps(capture), encoding="utf-8")
        ovpc.stop_collection()
    if initialized:
        ovpc.shutdown()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
