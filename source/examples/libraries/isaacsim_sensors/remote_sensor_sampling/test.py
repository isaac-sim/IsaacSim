# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify that the sensors sample the same values, bit for bit, in their own process as in the host's."""

from __future__ import annotations

import main as example
import numpy as np
from isaacsim.simulation import Period
from scene import CONTACT_OUTPUTS, IMU_OUTPUTS, RATE, RATE_HZ, TICKS

OUTPUTS = (*IMU_OUTPUTS, *CONTACT_OUTPUTS)
GRAVITY = 9.81  # m/s^2
WEIGHT = 1.0 * GRAVITY  # N, of the 1 kg cube
# At rest the solver settles near the weight; the falling cube reads almost no specific force.
REST_TOLERANCE = 0.15
FREE_FALL_LIMIT = 0.05  # m/s^2
# The cube falls 1 m, about 0.45 s, before it lands.
LANDING_WINDOW = (0.40, 0.55)  # s
PERIOD = Period(RATE)


def values(tick: example.Tick, name: str) -> np.ndarray:
    """Return the values of one output's frame in a tick, flattened."""
    frame = tick.frames[name]
    return np.frombuffer(frame.data, dtype=frame.dtype).astype(np.float64)


def check_cadence(ticks: list[example.Tick], sensor_rate_hz: int, mode: str) -> None:
    """Check when the outputs have new frames: none at time zero, then one on each due tick, held between.

    Args:
        ticks: The frames of one run.
        sensor_rate_hz: Rate at which the sensors sampled in that run.
        mode: ``local`` or ``remote``, for the messages.

    Raises:
        RuntimeError: Anything published at time zero or before the first due tick, no valid frame on a due tick, a
            due tick without a new frame or at another time, or a tick between samples with another frame.
    """
    every = RATE_HZ // sensor_rate_hz
    for name in OUTPUTS:
        if ticks[0].frames[name].status != "UNPUBLISHED":
            raise RuntimeError(f"{mode} {sensor_rate_hz} Hz: {name} has a frame at time zero.")
        for index in range(1, TICKS + 1):
            frame, previous = ticks[index].frames[name], ticks[index - 1].frames[name]
            if index < every:
                if frame.status != "UNPUBLISHED":
                    raise RuntimeError(f"{mode} {sensor_rate_hz} Hz: {name} has a frame before its first due tick.")
            elif index % every == 0:
                if frame.status != "VALID":
                    # Without a first frame in the remote mode, the likely cause is that the sensor process could not
                    # create its sensors, which it first tries in its slot's initialization activation.
                    cause = ""
                    if mode == "remote" and index == every:
                        cause = (
                            " Check initialization (sensor creation in the remote slot) in the sensor process's"
                            " warnings, or a sensor rate that differs from the host's."
                        )
                    raise RuntimeError(
                        f"{mode} {sensor_rate_hz} Hz: {name} has no valid frame at {ticks[index].time_ns} ns.{cause}"
                    )
                if index > every and frame.frame_id == previous.frame_id:
                    raise RuntimeError(f"{mode} {sensor_rate_hz} Hz: {name} has no new frame at tick {index}.")
                if frame.end_time != PERIOD.time_at(index):
                    raise RuntimeError(
                        f"{mode} {sensor_rate_hz} Hz: {name} at tick {index} ends at {frame.end_time} ns, "
                        f"not {PERIOD.time_at(index)} ns."
                    )
            elif frame != previous:
                raise RuntimeError(f"{mode} {sensor_rate_hz} Hz: {name} changed between samples at tick {index}.")


def check_equal(expected: list[example.Tick], actual: list[example.Tick], what: str) -> None:
    """Check that two runs read the same frames on every tick: status, ID, times, type, shape and bytes.

    Args:
        expected: The frames of the first run.
        actual: The frames of the second run.
        what: The comparison, for the messages.

    Raises:
        RuntimeError: The runs differ; the message names the first tick, output and field that differ.
    """
    if len(expected) != len(actual):
        raise RuntimeError(f"{what}: {len(expected)} ticks against {len(actual)}.")
    for index, (left, right) in enumerate(zip(expected, actual, strict=True)):
        for name in OUTPUTS:
            a, b = left.frames[name], right.frames[name]
            for field in ("status", "frame_id", "start_time", "end_time", "dtype", "shape", "data"):
                if getattr(a, field) != getattr(b, field):
                    detail = ""
                    if field == "data":
                        detail = f": {values(left, name)} against {values(right, name)}"
                    raise RuntimeError(f"{what}: tick {index}, {name}: the {field} differs{detail}.")


def check_physics(ticks: list[example.Tick], sensor_rate_hz: int) -> None:
    """Check that the samples show the fall, the landing and the rest, so the comparison is not of empty frames.

    Args:
        ticks: The frames of one run.
        sensor_rate_hz: Rate at which the sensors sampled in that run.

    Raises:
        RuntimeError: A sample holds a value that is not finite, the first sample is not of a free, spinning cube,
            contact does not begin at the landing, or the last sample is not of the cube at rest.
    """
    # The tolerances below, and the comparison of bytes, would pass NaN.
    for tick in ticks:
        for name in OUTPUTS:
            if tick.frames[name].status == "VALID" and not np.isfinite(values(tick, name)).all():
                raise RuntimeError(f"{sensor_rate_hz} Hz: {name} at {tick.time_ns} ns is {values(tick, name)}.")
    every = RATE_HZ // sensor_rate_hz
    first = ticks[every]
    if values(first, "InContact")[0] != 0 or values(first, "ForceMagnitude")[0] != 0:
        raise RuntimeError(f"{sensor_rate_hz} Hz: the cube is in contact in its first sample.")
    if abs(values(first, "SpecificForce")[2]) >= FREE_FALL_LIMIT:
        raise RuntimeError(f"{sensor_rate_hz} Hz: the falling cube reads {values(first, 'SpecificForce')} m/s^2.")
    if np.linalg.norm(values(first, "AngularVelocity")) <= 1.0:
        raise RuntimeError(f"{sensor_rate_hz} Hz: the cube does not spin: {values(first, 'AngularVelocity')} rad/s.")
    landing = next((tick.time_ns / 1e9 for tick in ticks[every:] if values(tick, "InContact")[0] != 0), None)
    if landing is None or not LANDING_WINDOW[0] <= landing <= LANDING_WINDOW[1]:
        raise RuntimeError(f"{sensor_rate_hz} Hz: contact begins at {landing} s, not within {LANDING_WINDOW} s.")
    last = ticks[-1]
    if abs(values(last, "ForceMagnitude")[0] - WEIGHT) > REST_TOLERANCE * WEIGHT:
        raise RuntimeError(f"{sensor_rate_hz} Hz: the force at rest is {values(last, 'ForceMagnitude')} N.")
    if abs(values(last, "SpecificForce")[2] - GRAVITY) > REST_TOLERANCE * GRAVITY:
        raise RuntimeError(f"{sensor_rate_hz} Hz: the cube at rest reads {values(last, 'SpecificForce')} m/s^2.")


def check_lag_detected(remote: list[example.Tick], local_60: list[example.Tick], sensor_rate_hz: int) -> int:
    """Check that the comparison would see a sample read one physics step late.

    Compares each due sample's values with the in-process 60 Hz run's values one physics step earlier.

    Args:
        remote: The frames of a remote run.
        local_60: The frames of the in-process run at 60 Hz, which has a sample after every physics step.
        sensor_rate_hz: Rate at which the sensors sampled in the remote run.

    Returns:
        The number of due ticks whose values differ from the previous step's.

    Raises:
        RuntimeError: No due tick differs, so a one-step-stale read would pass the comparison.
    """
    every = RATE_HZ // sensor_rate_hz
    due = range(max(2, every), TICKS + 1, every)
    differing = sum(
        any(remote[index].frames[name].data != local_60[index - 1].frames[name].data for name in OUTPUTS)
        for index in due
    )
    if differing == 0:
        raise RuntimeError(f"{sensor_rate_hz} Hz: samples one physics step apart are equal, so a stale read passes.")
    return differing


def main() -> None:
    """Run the example in process and remotely at 60 and 30 Hz, compare the runs, and check what they sampled.

    Raises:
        RuntimeError: A check failed.
    """
    runs = {}
    for sensor_rate_hz in (60, 30):
        local = runs["local", sensor_rate_hz] = example.main(sensor_rate_hz, in_process=True)
        remote = runs["remote", sensor_rate_hz] = example.main(sensor_rate_hz)
        check_cadence(local, sensor_rate_hz, "local")
        check_cadence(remote, sensor_rate_hz, "remote")
        check_equal(local, remote, f"{sensor_rate_hz} Hz, in process against remote")
        check_physics(local, sensor_rate_hz)
        differing = check_lag_detected(remote, runs["local", 60], sensor_rate_hz)
        print(
            f"At {sensor_rate_hz} Hz the remote sensors sampled the same {TICKS} ticks as in process, bit for bit; "
            f"{differing} samples differ from the previous physics step."
        )
    # Runs in one process leave nothing behind that changes a later run.
    check_equal(runs["remote", 60], example.main(60), "60 Hz, first remote run against a later one")
    print("Remote sensor sampling test passed.")


if __name__ == "__main__":
    main()
