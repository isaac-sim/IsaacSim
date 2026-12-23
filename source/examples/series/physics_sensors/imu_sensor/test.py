# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check that the IMU reads no specific force in free fall and the ground's push of 9.81 m/s^2 upward at rest."""

from __future__ import annotations

from unittest.mock import patch

import main as example
import numpy as np

# How far a reading may be from the ideal value, in m/s^2, within what the engine's integrator and contacts settle to.
TOLERANCE = 0.1
STANDARD_GRAVITY = 9.81


def main() -> None:
    """Run the example and check the specific force of the samples that it reports.

    Raises:
        RuntimeError: A phase was not reported, the cube does not read zero in free fall, or it does not read +9.81
            m/s^2 along its z axis at rest.
    """
    with patch.object(example, "_print_sample") as print_sample:
        example.main()
    # Each report passes its phase label, its time and its sample.
    samples = {call.args[0]: call.args[2] for call in print_sample.call_args_list}
    for label in ("Free fall", "At rest"):
        if label not in samples:
            raise RuntimeError(f"The example reported no {label!r} sample.")

    # In free fall the body accelerates with gravity, so the accelerometer feels nothing.
    free_fall = samples["Free fall"].specific_force.numpy()
    if np.linalg.norm(free_fall) > TOLERANCE:
        raise RuntimeError(f"In free fall the IMU read a specific force of {free_fall} m/s^2, not zero.")
    # At rest the ground pushes up against gravity. The cube spins about its z axis and lands flat, so its z axis is up.
    at_rest = samples["At rest"].specific_force.numpy()
    if not np.allclose(at_rest, [0.0, 0.0, STANDARD_GRAVITY], atol=TOLERANCE):
        raise RuntimeError(f"At rest the IMU read a specific force of {at_rest} m/s^2, not 9.81 m/s^2 up.")
    print("The IMU read no specific force in free fall and 9.81 m/s^2 upward at rest.")


if __name__ == "__main__":
    main()
