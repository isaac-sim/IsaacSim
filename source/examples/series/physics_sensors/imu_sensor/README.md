<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Measure rigid-body motion with the IMU model

`main.py` drops a spinning cube and measures it with the ideal IMU model, `ImuModel` from
`isaacsim.sensors.models`. It reports the orientation, angular velocity, specific force, and
coordinate acceleration in free fall and at rest.

After each physics step the example reads the body's world orientation, angular velocity, and
linear acceleration from `RigidBody` and passes them to `ImuModel.measure()`. The model is the C++
model that the built-in IMU sensor uses. It is ideal: it has no noise, bias, latency, or filter, and
it sits at the origin of the body with the axes of the body. The engine's acceleration includes
gravity, so the specific force reads about zero in free fall and +9.81 m/s^2 upward at rest.
`test.py` runs the example and checks both readings.
