<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Physics sensors

These examples measure a falling body with the ideal IMU model and read the joint state of a
simulated articulation into a joint state sample. Both come from `isaacsim.sensors.models`;
the physics state comes from `RigidBody` and `Articulation` in `isaacsim.client.prims.physics` over a
finalized `LocalContext`.
