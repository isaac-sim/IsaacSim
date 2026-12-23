# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Benchmark one physics sensor through the sensor participant, and time each phase of every frame.

With ``--sensor all`` or ``--engine all``, run each combination in turn and print one table of their phases.
"""

from __future__ import annotations

import argparse
import json
import os
import tempfile
import uuid
from pathlib import Path

# Python libraries decide at import which modes their profiling regions keep, so select them before any import: record
# durations for the phase report, and emit NVTX ranges for an Nsight trace.
import ovperf_collector as ovpc

ovpc.configure(modes=ovpc.InstrumentationMode.NVTX | ovpc.InstrumentationMode.RECORD)

DEFAULT_OUTPUT_DIR = Path(
    os.environ.get("ISAACSIM_BENCHMARK_OUTPUT_DIR") or Path(tempfile.gettempdir()) / "isaacsim-benchmarks"
).expanduser()


def main() -> None:
    """Run the workload, then report the phases of its measured frames.

    Raises:
        RuntimeError: The benchmark result reports an invalid status.
    """
    # Imported after the collector is configured.
    from isaacsim.performance.benchmarking import benchmark
    from matrix import run_matrix, run_name
    from phases import FRAME_REGION, format_report, split_frames
    from workload import DEVICES, ENGINES, MODES, PLACEMENTS, SENSORS, Workload

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sensor", choices=(*SENSORS, "all"), default="imu", help="all: run every sensor")
    parser.add_argument("--engine", choices=(*ENGINES, "all"), default="physx", help="all: run every engine")
    parser.add_argument("--physics-device", choices=DEVICES, default="cpu")
    parser.add_argument("--mode", choices=MODES, default="full", help="physics only, add sensors, or also read them")
    parser.add_argument(
        "--placement",
        choices=PLACEMENTS,
        default="in-process",
        help="remote: run the sensors in a process of their own",
    )
    parser.add_argument("--time-step", type=float, default=0.005, help="physics step and simulated time per frame (s)")
    parser.add_argument("--sensor-rate", type=float, default=0.0, help="sensor rate in Hz; 0 uses the physics rate")
    parser.add_argument("--warmup-frames", type=int, default=100)
    parser.add_argument("--measured-frames", "--num-frames", type=int, default=1000)
    parser.add_argument(
        "--output",
        type=Path,
        help="result JSON; the phase report is saved beside it as *.phases.json. With all: the results directory",
    )
    parser.add_argument(
        "--capture-collector",
        action="store_true",
        help="save the collector capture and report the phases of each frame",
    )
    parser.add_argument("--benchmark-id", help="Result ID for a single in-process benchmark case")
    args = parser.parse_args()
    if args.benchmark_id and (args.placement == "remote" or "all" in (args.sensor, args.engine)):
        parser.error("--benchmark-id requires one in-process sensor and engine")
    if args.placement == "remote" and args.mode == "physics":
        parser.error("--placement remote needs the sensors: --mode sensors or full")

    if "all" in (args.sensor, args.engine):
        # The other options apply to every run, which always captures the collector.
        arguments = [
            f"--physics-device={args.physics_device}",
            f"--mode={args.mode}",
            f"--placement={args.placement}",
            f"--time-step={args.time_step}",
            f"--sensor-rate={args.sensor_rate}",
            f"--warmup-frames={args.warmup_frames}",
            f"--measured-frames={args.measured_frames}",
        ]
        sensors = SENSORS if args.sensor == "all" else (args.sensor,)
        engines = ENGINES if args.engine == "all" else (args.engine,)
        print(run_matrix(sensors, engines, args.output or DEFAULT_OUTPUT_DIR, arguments, args.placement))
        return

    parameters = {
        "sensor": args.sensor,
        "engine": args.engine,
        "physics_device": args.physics_device,
        "mode": args.mode,
        "time_step": args.time_step,
        "sensor_rate": args.sensor_rate,
        "placement": args.placement,
    }
    # The remote placement measures another workload, so its results have their own ID.
    remote = args.placement == "remote"
    workflow = benchmark.workflow(
        "benchmarks.sensors.physics.remote" if remote else args.benchmark_id or "benchmarks.sensors.physics",
        metrics=("simulation",),
        simulated_time="time_step",
        warmup_frames=args.warmup_frames,
        measured_frames=args.measured_frames,
        completion="fetched",
        resources=("cpu", "gpu"),
    )(Workload)
    # The result always has a known path, because the phase report reads the collector capture saved beside it.
    output = args.output or DEFAULT_OUTPUT_DIR / f"{run_name(args.sensor, args.engine, args.placement)}_result.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    if remote and args.capture_collector:
        # The sensor process records its own regions under a name of this run's; the phase report adds them to this
        # process's.
        Workload.remote_capture = output.with_name(f"{output.stem}.{uuid.uuid4().hex}.remote.json")
    result = benchmark.run(workflow, parameters=parameters, output=output, capture_collector=args.capture_collector)
    if not result["status"]["valid"]:
        raise RuntimeError(result["status"]["errors"])
    if args.capture_collector:
        report = split_frames(output, FRAME_REGION)
        report_path = output.with_name(f"{output.stem}.phases.json")
        report_path.write_text(json.dumps(report, indent=2, sort_keys=True), encoding="utf-8")
        print(format_report(report))
        print(f"Phases: {report_path}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
