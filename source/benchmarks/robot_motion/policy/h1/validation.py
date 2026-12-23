# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate forward walking from timestamped policy observations."""

from __future__ import annotations

import math
from collections.abc import Sequence


def validate_walking_speed(ticks: Sequence[int], positions: Sequence[float], physics_dt: float, command: float) -> None:
    """Require settled forward speed within 30 percent of the positive command.

    The second half of the observations excludes the initial transient. Sample
    tick differences, rather than sample count, determine the simulated duration.
    The tolerance matches the H1 locomotion example's command-tracking check.

    Args:
        ticks: Physics tick associated with each root-position observation.
        positions: Forward root positions in meters, ordered with the ticks.
        physics_dt: Simulated seconds per physics tick.
        command: Positive forward speed command in meters per second.

    Raises:
        RuntimeError: The command or timestep is invalid, the settled window is
            too short, or the observed speed does not track the command.

    Example:

        .. code-block:: python

            from validation import validate_walking_speed

            validate_walking_speed([0, 4, 8, 12], [0.0, 0.01, 0.02, 0.03], 0.005, 0.5)
    """
    if not (math.isfinite(command) and command > 0 and math.isfinite(physics_dt) and physics_dt > 0):
        raise RuntimeError("Walking validation requires a positive finite command and physics timestep.")
    if len(ticks) != len(positions) or len(ticks) < 4:
        raise RuntimeError("Walking validation needs at least four timestamped policy poses.")
    settled = len(ticks) // 2
    elapsed = (ticks[-1] - ticks[settled]) * physics_dt
    if elapsed <= 0:
        raise RuntimeError("Walking validation needs a positive settled observation duration.")
    speed = float(positions[-1] - positions[settled]) / elapsed
    if not math.isfinite(speed) or abs(speed - command) >= 0.3 * command:
        raise RuntimeError(f"Settled forward speed {speed:.3f} m/s does not track the {command:g} m/s command.")
