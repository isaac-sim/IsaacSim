# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run several sensor and engine combinations, and tabulate their phases side by side."""

from __future__ import annotations

import json
import subprocess
import sys
from collections.abc import Sequence
from pathlib import Path

import numpy as np
from phases import FRAME_REGION, frame_samples

STEP = "Simulation.step"
SENSOR = "SensorParticipant.executeNative"
SEAL = "WorldState.advanceWriteFloor"
PHYSICS = {
    "physx": (
        "OvPhysxAdapter._doSimulate",
        "OvPhysxAdapter._doFetchResults",
        "OvPhysxAdapter._doPublishTransformsAt.publish",
    ),
    "newton": ("NewtonStage.step", "_BodyPoses.write"),
}

# The regions that time each engine's solve and its write of the body poses, and each sensor's engine read and model.
SOLVE = {"physx": "OvPhysxAdapter._doSimulate", "newton": "NewtonStage.step"}
POSE_WRITE = {"physx": "OvPhysxAdapter._doPublishTransformsAt.publish", "newton": "_BodyPoses.write"}
ENGINE_READ = {
    "imu": "ImuSensor.readSampleState",
    "joint_state": "JointStateSensor.readJointState",
    "contact": "ContactSensor.readForceMagnitude",
}
MODEL = {"imu": "ImuSensor.compute.model"}
SENSOR_WRITE = "SensorParticipant._publishAll.write"
GAPS = ("Before physics (untimed)", "Physics to sensors (untimed)", "After sensors (untimed)")


def run_name(sensor: str, engine: str, placement: str = "in-process") -> str:
    """Return the name that a combination's files start with.

    Args:
        sensor: The sensor of the combination.
        engine: The engine of the combination.
        placement: Where the sensor participant runs.

    Returns:
        The name, which ends in ``_remote`` for the remote placement.
    """
    return f"physics_sensors_{sensor}_{engine}" + ("_remote" if placement == "remote" else "")


def result_path(directory: Path, sensor: str, engine: str, placement: str = "in-process") -> Path:
    """Return where a combination's result is saved.

    Args:
        directory: The directory of the results.
        sensor: The sensor of the combination.
        engine: The engine of the combination.
        placement: Where the sensor participant runs.

    Returns:
        The result JSON path.
    """
    return directory / f"{run_name(sensor, engine, placement)}_result.json"


def _covered_time(window: tuple[float, float], spans: Sequence[tuple[float, float]]) -> float:
    """Return seconds covered by the union of spans clipped to a window."""
    cursor = window[0]
    covered = 0.0
    for start, end in sorted(spans):
        start, end = max(start, cursor), min(end, window[1])
        if end > start:
            covered += end - start
            cursor = end
    return covered


def _untimed(result: Path, engine: str) -> list[float | None]:
    """Return per-frame gap medians and their recorded seal breakdowns in milliseconds.

    Args:
        result: A result saved with its collector capture.
        engine: The engine of the run.

    Returns:
        The median of each window of :data:`GAPS`, in order, then of the physics time between its timed regions, and
        of the frame's time outside the step and the host read. Then the seal and remaining overhead medians
        for each gap. Missing seal records produce None for those breakdowns. Empty if no frame ran both participants.
    """
    frames, samples = frame_samples(result, FRAME_REGION)
    parts = []
    for (frame_start, frame_end, _), frame in zip(frames, samples, strict=True):

        def spans(names: Sequence[str], frame: list = frame) -> list[tuple[float, float]]:
            return [(start, end) for name, start, end, _ in frame if name in names]

        steps, physics, sensor = spans((STEP,)), spans(PHYSICS[engine]), spans((SENSOR,))
        if len(steps) != 1 or not physics or len(sensor) != 1:
            continue
        windows = [
            (steps[0][0], min(start for start, _ in physics)),
            (max(end for _, end in physics), sensor[0][0]),
            (sensor[0][1], steps[0][1]),
        ]
        seals = spans((SEAL,))
        breakdown = []
        for window in windows:
            seal_time = _covered_time(window, seals)
            breakdown.extend((seal_time, window[1] - window[0] - seal_time) if seals else (None, None))
        timed_physics = sum(end - start for start, end in spans((SOLVE[engine], POSE_WRITE[engine])))
        step = steps[0][1] - steps[0][0]
        read = sum(end - start for start, end in spans(("Simulation.readAttributes",)))
        parts.append(
            [end - start for start, end in windows]
            + [windows[1][0] - windows[0][1] - timed_physics, frame_end - frame_start - step - read]
            + breakdown
        )
    return [
        None if any(value is None for value in column) else float(np.median(column)) * 1e3
        for column in zip(*parts, strict=True)
    ]


def tabulate(results: Path, sensors: Sequence[str], engines: Sequence[str], placement: str = "in-process") -> str:
    """Tabulate the median per-frame phases of saved results as a Markdown table, one column per combination.

    The rows follow a frame in time, after the frame total: the step waits before physics, physics solves and writes
    the poses, the step hands over to the sensor participant, which reads the engine, runs the model, and writes the
    sample, the step returns, and the benchmark reads the output on the host. The top-level rows cover the whole frame,
    and the rows under a row cover it, so each adds up to its total; medians add up only approximately. Each untimed
    row is a gap between the main participant regions. Its seal time is measured from the same capture,
    clipping seal spans to that gap. Remaining overhead is computed per frame before taking its median; it can
    include scheduling and other work outside the recorded regions, and in remote runs the transport between the
    processes, which its label then names.

    The table is plain ASCII, so that any console can print it: a part of a phase starts with ``-``, and ``n/a`` marks
    a value that the combination does not have.

    Args:
        results: The directory of the results, saved with their collector captures.
        sensors: The sensors to tabulate.
        engines: The engines to tabulate.
        placement: Where the sensor participant ran, which selects the results' file names.

    Returns:
        The table.
    """
    columns = [(engine, sensor) for engine in engines for sensor in sensors]
    # In remote runs, what the stage seals leave of a gap also holds the transport between the processes.
    rest_label = "- transport and remaining overhead" if placement == "remote" else "- remaining overhead"
    # Row labels in order, and each row's values; labels repeat, so rows are kept by position.
    labels: list[str] = []
    values: list[list[str]] = []

    def add(row: int, label: str, index: int, value: float | None) -> int:
        if row == len(labels):
            labels.append(label)
            values.append(["n/a"] * len(columns))
        values[row][index] = "n/a" if value is None else f"{value:.2f}"
        return row + 1

    for index, (engine, sensor) in enumerate(columns):
        path = result_path(results, sensor, engine, placement)
        phases = json.loads(path.with_name(f"{path.stem}.phases.json").read_text(encoding="utf-8"))["phases"]

        def median(name: str | None) -> float | None:
            return phases[name]["p50_ms"] if name in phases else None

        gaps = _untimed(path, engine) or [None] * (len(GAPS) * 3 + 2)

        def gap(row: int, window: int) -> int:
            row = add(row, GAPS[window], index, gaps[window])
            offset = len(GAPS) + 2 + window * 2
            row = add(row, "- stage seals", index, gaps[offset])
            return add(row, rest_label, index, gaps[offset + 1])

        row = add(0, "**Frame**", index, median(FRAME_REGION))
        row = gap(row, 0)
        row = add(row, "Physics solve", index, median(SOLVE[engine]))
        row = add(row, "Physics pose write", index, median(POSE_WRITE[engine]))
        row = add(row, "Physics, other", index, gaps[len(GAPS)])
        row = gap(row, 1)
        participant = median(SENSOR)
        sensor_parts = [median(ENGINE_READ[sensor]), median(MODEL.get(sensor)), median(SENSOR_WRITE)]
        row = add(row, "Sensor participant", index, participant)
        row = add(row, "- engine read", index, sensor_parts[0])
        row = add(row, "- IMU model", index, sensor_parts[1])
        row = add(row, "- stage write", index, sensor_parts[2])
        # The participant's work between its timed parts: mapping, fetching, and preparing the outputs.
        other = None if participant is None else participant - sum(part or 0.0 for part in sensor_parts)
        row = add(row, "- other", index, other)
        row = gap(row, 2)
        row = add(row, "Host read of the output", index, median("Simulation.readAttributes"))
        add(row, "Outside the step (untimed)", index, gaps[len(GAPS) + 1])
    # Newton computes the joint forces that the joint state sensor reports only on request, which adds solver work.
    flagged = [(engine, sensor) == ("newton", "joint_state") for engine, sensor in columns]
    header = (
        "| | " + " | ".join(f"{e} {s}" + ("*" if f else "") for (e, s), f in zip(columns, flagged, strict=True)) + " |"
    )
    lines = [header, "|---" * (len(columns) + 1) + "|"]
    lines += [f"| {label} | " + " | ".join(row) + " |" for label, row in zip(labels, values, strict=True)]
    if any(flagged):
        lines += ["", "\\* Newton computes the joint forces for the Efforts output (`link_incoming_joint_force`)."]
    return "\n".join(lines)


def run_matrix(
    sensors: Sequence[str],
    engines: Sequence[str],
    directory: Path,
    arguments: Sequence[str],
    placement: str = "in-process",
) -> str:
    """Run each combination in its own process with the collector capture, then tabulate the results.

    Args:
        sensors: The sensors to run.
        engines: The engines to run.
        directory: The directory of the results.
        arguments: The other benchmark options, passed to every run.
        placement: Where the sensor participant runs; ``arguments`` also pass it to every run.

    Returns:
        The table.
    """
    directory.mkdir(parents=True, exist_ok=True)
    for engine in engines:
        for sensor in sensors:
            # One process per run: an engine and its stage are set up once per process.
            subprocess.run(
                [
                    sys.executable,
                    str(Path(__file__).with_name("main.py")),
                    "--sensor",
                    sensor,
                    "--engine",
                    engine,
                    "--output",
                    str(result_path(directory, sensor, engine, placement)),
                    "--capture-collector",
                    *arguments,
                ],
                check=True,
            )
    table = tabulate(directory, sensors, engines, placement)
    table_name = "physics_sensors_remote_table.md" if placement == "remote" else "physics_sensors_table.md"
    (directory / table_name).write_text(table + "\n", encoding="utf-8")
    return table
