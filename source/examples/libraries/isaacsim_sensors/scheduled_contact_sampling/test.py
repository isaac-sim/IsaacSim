# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify that the contact sensor reports the cube's landing in the samples that the example reports."""

from __future__ import annotations

import argparse
import subprocess
import sys
from unittest.mock import patch

import main as example
import numpy as np
from isaacsim.context.local import LocalContext
from isaacsim.sensors.outputs import OutputFrames, OutputSelection

# The cube rests on the ground, which pushes up with its weight, within what the engines' solvers settle to.
WEIGHT = example.CUBE_MASS * 9.81  # N
TOLERANCE = 0.15


def run(engine: str, sensor_rate_hz: float) -> None:
    """Run the example and check that the cube starts free, then rests on the ground with its weight.

    Args:
        engine: Physics engine used by the example.
        sensor_rate_hz: Rate at which the sensor samples.

    Raises:
        RuntimeError: A report has no sample, the cube is in contact in the first report, never touches the ground, or
            the force or the impulse at rest is not the cube's weight.
    """
    forces: list[float] = []
    contact_heights: list[float] = []
    impulses: list[float] = []
    read_output_frames = example.read_output_frames

    def record_frames(context: LocalContext, selections: list[OutputSelection]) -> OutputFrames:
        """Record the force and the contact heights as the example reads them for display."""
        result = read_output_frames(context, selections)
        if all(frame.valid for frame in result.frames):
            # Each RenderVar is named after the output it publishes.
            by_source = {frame.path.rsplit("/", 1)[-1]: frame for frame in result.frames}
            forces.append(float(by_source["ForceMagnitude"].field().numpy().reshape(-1)[0]))
            contacts = by_source["Contacts"].field().numpy().reshape(-1, len(example.CONTACT_CHANNELS), 3)
            contact_heights.extend(float(position[2]) for position, _ in contacts)
            # The impulses add up to the cube's weight times the physics step, whatever the sensor's own rate.
            impulses.append(float(sum(impulse[2] for _, impulse in contacts)))
        return result

    with patch.object(example, "read_output_frames", record_frames):
        example.main(engine, sensor_rate_hz)

    if len(forces) != example.REPORTS:
        raise RuntimeError(f"Expected {example.REPORTS} force samples, got {len(forces)}.")
    if forces[0] != 0.0:
        raise RuntimeError("The cube was in contact in the first report, before it landed.")
    if min(forces[-3:]) <= 0.0:
        raise RuntimeError("The sensor stopped reporting contact while the cube rested on the ground.")
    if max(forces) <= 0.0 or not contact_heights:
        raise RuntimeError("The sensor reported no contact after the cube landed.")
    # The cube rests on the ground plane, so its contact points are at the height of the plane.
    if not np.allclose(contact_heights, 0.0, atol=0.05):
        raise RuntimeError(f"The contacts are not on the ground: heights {contact_heights}.")
    # At rest, the force is the cube's weight, and the impulse of the physics step before the sample is that weight
    # times the step, not the time between the samples.
    if abs(forces[-1] - WEIGHT) > TOLERANCE * WEIGHT:
        raise RuntimeError(f"The force at rest is {forces[-1]} N, not the weight of {WEIGHT} N.")
    expected = WEIGHT / example.RATE_HZ
    if abs(impulses[-1] - expected) > TOLERANCE * expected:
        raise RuntimeError(f"The impulse at rest is {impulses[-1]} N*s, not {expected} N*s.")
    print(f"At {sensor_rate_hz} Hz, the sensor reported the cube's contact points, its weight and its impulse.")


def main(engine: str = example.DEFAULT_ENGINE) -> None:
    """Check the example with the sensor at the physics rate and at half of it.

    Args:
        engine: Physics engine used by the example.

    Raises:
        RuntimeError: The Newton process fails, reports leaks or omits the expected sample summary.
    """
    if engine == "newton":
        # Binding diagnostics appear only when the interpreter exits. Exercise the standalone example as well.
        result = subprocess.run(
            [sys.executable, example.__file__, "--engine", engine],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=720,
        )
        print(result.stdout, end="")
        if (
            result.returncode
            or "nanobind: leaked" in result.stdout
            or "Read 8 valid contact samples." not in result.stdout
        ):
            raise RuntimeError(
                f"Newton contact example failed to run and shut down cleanly (exit {result.returncode})."
            )

    for sensor_rate_hz in (example.RATE_HZ, example.RATE_HZ / 2):
        run(engine, sensor_rate_hz)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--engine", choices=example.ENGINES, default=example.DEFAULT_ENGINE)
    arguments = parser.parse_args()
    main(arguments.engine)
