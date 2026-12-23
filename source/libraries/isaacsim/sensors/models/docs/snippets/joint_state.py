# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check that a joint state sample can be used before reading it."""

# [start-joint-state]
import warp as wp
from isaacsim.sensors.models import JointStateSample

positions = wp.array([0.5, 0.1], dtype=wp.float64)  # one value for each DOF, in radians or meters
velocities = wp.array([1.0, float("nan")], dtype=wp.float64)
state = JointStateSample(positions, velocities)  # no efforts: the engine serves no projected joint forces
# state.is_usable(2) is False: a velocity is not finite.
# [end-joint-state]

assert state.efforts is None
assert not state.is_usable(2)
assert JointStateSample(positions, positions).is_usable(2)
