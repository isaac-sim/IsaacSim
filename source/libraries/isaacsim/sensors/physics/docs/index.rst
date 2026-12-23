.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-sensors-physics-library:

isaacsim-sensors-physics
========================

Use ``isaacsim-sensors-physics`` to simulate sensors from body and articulation data. The library
reads the data through ``isaacsim.client``, applies the measurement models in
``isaacsim.sensors.models``, and makes the sensors available through an OVSensors provider. Your
application manages the physics engine and simulation schedule.

The distribution has two modules:

* :ref:`isaacsim-sensors-physics-sensor` implements the IMU, noisy IMU, joint state and contact
  sensor models, and ``makePhysicsProvider``, which creates the physics provider that a sensor
  participant runs. There is no raycast sensor model, so nothing serves an ``IsaacRaycastSensor``.
* :ref:`isaacsim-sensors-physics-providers` serves those sensors over a simulation data context.

The separate ``isaacsim-sensors-models`` package supplies the ideal/noisy IMU mathematics and
filtering. ``isaacsim-sensors-interfaces`` supplies the shared contracts. The
``isaacsim-sensors-participant`` package schedules providers and publishes their samples.

The physics package builds when a complete OVSensors package is available.
