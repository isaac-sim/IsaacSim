# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run each sensor for a few frames in both placements, and check their results and that they sample the same frames."""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

# A region that each sensor's frames must contain, beside the sensor participant's own.
SENSOR_REGIONS = {
    "imu": "ImuSensor.readSampleState",
    "joint_state": "JointStateSensor.readJointState",
    "contact": "ContactSensor.readForceMagnitude",
}
PARTICIPANT_REGION = "SensorParticipant.executeNative"
MEASURED_FRAMES = 20
# Frames that each placement samples for the comparison, after the benchmark's setup.
COMPARED_FRAMES = 10


def _run_checked(command: list[str]) -> None:
    """Check the process through shutdown, when nanobind can report leaks even on a successful exit.

    Args:
        command: The benchmark or frame sampling command.

    Raises:
        AssertionError: A process reports leaked bindings.
        subprocess.CalledProcessError: A process exits with a nonzero status.
    """
    marker = b"nanobind: leaked"
    tail = b""
    leaked = False
    # Forward diagnostics as they arrive so the runner retains them if it times out the process tree.
    with subprocess.Popen(command, stderr=subprocess.PIPE) as process:
        assert process.stderr is not None
        while chunk := process.stderr.read1():
            sys.stderr.buffer.write(chunk)
            sys.stderr.buffer.flush()
            # The marker can span two reads, even when the process writes one line.
            data = tail + chunk
            leaked = leaked or marker in data
            tail = data[-len(marker) :]
        if status := process.wait():
            raise subprocess.CalledProcessError(status, command)
    if leaked:
        raise AssertionError(f"Leaked bindings at shutdown: {command}")


def sample_frames(sensor: str, engine: str, placement: str, output: Path) -> None:
    """Run the workload for a few frames and save every output's frame after each, with its values as hex.

    Args:
        sensor: The sensor to run.
        engine: The engine to run.
        placement: Where the sensor participant runs.
        output: The JSON file to write.

    Raises:
        AssertionError: A remote run has no sensor process of its own.
    """
    from isaacsim.sensors.outputs import read_output_frames
    from workload import Workload

    workload = Workload(sensor=sensor, engine=engine, placement=placement)
    frames = []
    try:
        workload.setup()
        if placement == "remote" and (workload.child is None or workload.child.poll() is not None):
            raise AssertionError("the remote run has no running sensor process")
        for _ in range(COMPARED_FRAMES):
            workload.simulation.step(
                workload.period.time_at(workload.frames + 1) - workload.period.time_at(workload.frames)
            )
            workload.frames += 1
            frames.append(
                [
                    {
                        "status": frame.status.name,
                        "frame_id": frame.frame_id,
                        "start_time": frame.start_time,
                        "end_time": frame.end_time,
                        "values": frame.field().numpy().tobytes().hex() if frame.valid else None,
                        "dtype": str(frame.field().numpy().dtype) if frame.valid else None,
                        "shape": list(frame.field().numpy().shape) if frame.valid else None,
                    }
                    for frame in read_output_frames(workload.context, workload.selections).frames
                ]
            )
    finally:
        workload.teardown()
    output.write_text(json.dumps(frames), encoding="utf-8")


def check_placements_agree(engine: str, directory: Path) -> None:
    """Sample every sensor in each placement, each in its own process, and require the same frames, bit for bit.

    Args:
        engine: The engine to run.
        directory: Where to save the frames.

    Raises:
        AssertionError: The placements sample different frames, or a sensor has no valid frame to compare.
    """
    for sensor in SENSOR_REGIONS:
        runs = {}
        for placement in ("in-process", "remote"):
            path = directory / f"frames_{sensor}_{placement}.json"
            command = [sys.executable, __file__, "--engine", engine, "--sample", sensor, placement, str(path)]
            _run_checked(command)
            runs[placement] = json.loads(path.read_text(encoding="utf-8"))
        if not all(frame["values"] for frames in runs["in-process"] for frame in frames):
            raise AssertionError(f"{sensor}: an output has no valid frame to compare")
        for index, (local, remote) in enumerate(zip(runs["in-process"], runs["remote"], strict=True)):
            if local != remote:
                raise AssertionError(f"{sensor}: frame {index} differs: {local} in process, {remote} remote")


def check_matrix(engine: str, directory: Path, placement: str) -> None:
    """Run every sensor in one placement through the combination mode, and check the results and phase reports.

    A remote run also must not run the sensor participant in the benchmark's process: the benchmark's own capture has
    no participant region, and the regions that the phase report adds come from another process.

    Args:
        engine: The engine to run.
        directory: The results directory.
        placement: Where the sensor participant runs.

    Raises:
        AssertionError: A result is invalid, has the wrong sample count, or misses a sensor phase, a remote run's
            participant ran in the benchmark's process, or the table misses an untimed part of the frame or its seal
            breakdown, or a frame has no stage seal.
    """
    _run_checked(
        [
            sys.executable,
            str(Path(__file__).with_name("main.py")),
            "--sensor",
            "all",
            "--engine",
            engine,
            "--placement",
            placement,
            "--warmup-frames",
            "2",
            "--measured-frames",
            str(MEASURED_FRAMES),
            "--output",
            str(directory),
        ]
    )
    suffix = "_remote" if placement == "remote" else ""
    for sensor, region in SENSOR_REGIONS.items():
        output = directory / f"physics_sensors_{sensor}_{engine}{suffix}_result.json"
        result = json.loads(output.read_text(encoding="utf-8"))
        if not result["status"]["valid"]:
            raise AssertionError(f"{sensor} {placement}: {result['status']}")
        expected_id = "benchmarks.sensors.physics" + (".remote" if placement == "remote" else "")
        if result["benchmark"]["id"] != expected_id:
            raise AssertionError(f"{sensor} {placement}: the result ID is {result['benchmark']['id']}")
        if len(result["metrics"]["duration_ms"]["samples"]) != MEASURED_FRAMES:
            raise AssertionError(f"{sensor} {placement}: unexpected measured sample count")
        phases = json.loads(output.with_name(f"{output.stem}.phases.json").read_text(encoding="utf-8"))
        if phases["frames"] != MEASURED_FRAMES:
            raise AssertionError(f"{sensor} {placement}: the phase report covers {phases['frames']} frames")
        for name in (PARTICIPANT_REGION, region):
            if phases["phases"].get(name, {}).get("calls_per_frame") != [1]:
                raise AssertionError(f"{sensor} {placement}: {name} is not recorded once in every frame")
        seal_calls = phases["phases"].get("WorldState.advanceWriteFloor", {}).get("calls_per_frame", [])
        if not seal_calls or min(seal_calls) < 1:
            raise AssertionError(f"{sensor} {placement}: stage sealing is not recorded in every frame")
        if placement == "remote":
            capture = json.loads(output.with_name(result["environment"]["collector"]["artifact"]).read_text())["run"]
            name = capture["metadata"]["benchmarks.sensors.physics.remote_capture"]
            remote = json.loads(output.with_name(name).read_text(encoding="utf-8"))
            if (
                any(PARTICIPANT_REGION in entry["name"] for entry in capture["series"])
                or remote["pid"] == capture["pid"]
            ):
                raise AssertionError(f"{sensor} remote: the sensor participant ran in the benchmark's process")
    table_name = "physics_sensors_remote_table.md" if placement == "remote" else "physics_sensors_table.md"
    table = (directory / table_name).read_text(encoding="utf-8")
    untimed = [line for line in table.splitlines() if "(untimed)" in line]
    if len(untimed) != 4 or any("n/a" in line for line in untimed):
        raise AssertionError(f"the {placement} table misses an untimed part of the frame:\n{table}")
    rest = "- transport and remaining overhead" if placement == "remote" else "- remaining overhead"
    for label in ("- stage seals", rest):
        rows = [line for line in table.splitlines() if line.startswith(f"| {label} |")]
        if len(rows) != 3 or any("n/a" in line for line in rows):
            raise AssertionError(f"the {placement} table misses {label}:\n{table}")


def main() -> None:
    """Run every sensor on the chosen engine in both placements, check their results, and compare their frames."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--engine", choices=("physx", "newton"), default="physx")
    parser.add_argument("--sample", nargs=3, metavar=("SENSOR", "PLACEMENT", "OUTPUT"), help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.sample:
        sample_frames(args.sample[0], args.engine, args.sample[1], Path(args.sample[2]))
        return
    with tempfile.TemporaryDirectory() as directory:
        check_placements_agree(args.engine, Path(directory))
        for placement in ("in-process", "remote"):
            check_matrix(args.engine, Path(directory), placement)
    print("Benchmark smoke test passed.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
