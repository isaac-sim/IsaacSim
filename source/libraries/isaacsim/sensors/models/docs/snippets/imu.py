# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Measure the IMU sample of a rigid body turned a quarter turn about z."""

import numpy as np

# [start-imu]
import warp as wp
from isaacsim.sensors.models import ImuModel

imu = ImuModel(gravity=wp.array([0.0, 0.0, -9.81], dtype=wp.float64))
sample = imu.measure(
    orientation=wp.array([0.0, 0.0, 1.0, 1.0], dtype=wp.float64),  # body to world, (x, y, z, w), not normalized
    linear_acceleration=wp.array([1.0, 0.0, 0.0], dtype=wp.float64),  # world frame, with gravity, as engines report
    angular_velocity=wp.array([0.0, 0.0, 0.5], dtype=wp.float64),
)
# sample.specific_force.numpy() is [0.0, -1.0, 9.81]: the acceleration less gravity, in the body frame.
# [end-imu]

assert np.allclose(sample.specific_force.numpy(), [0.0, -1.0, 9.81]), sample.specific_force.numpy()
assert np.allclose(sample.coordinate_acceleration.numpy(), [0.0, -1.0, 0.0])
assert np.allclose(sample.angular_velocity.numpy(), [0.0, 0.0, 0.5])
assert np.allclose(sample.orientation.numpy(), [0.0, 0.0, np.sqrt(0.5), np.sqrt(0.5)])
