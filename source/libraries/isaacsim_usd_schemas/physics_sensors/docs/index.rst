.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-physics-sensor-schema-library:

==============================
isaacsim-physics-sensor-schema
==============================

Use this codeless schema package to describe contact, IMU, joint state, and physics
raycast sensors in USD assets without a simulator or rendering runtime.

.. literalinclude:: snippets/contact_sensor.py
   :language: python
   :start-after: # [start-define]
   :end-before: # [end-define]

Import the package before creating a stage or querying the USD schema registry.
The wheel includes the upstream OmniSensor schema resources needed by the physics
APIs. It does not include renderer binaries. Both Isaac Sim USD backends register
the physics schema resources automatically.

The Python import and OpenUSD adapter reject an already registered legacy sensor plugin.
Remove older sensor schema plugins, including versions bundled with older robot schema wheels,
and restart the process. Existing contact, IMU, and raycast USD assets remain supported;
they do not require the legacy plugin.

Define physics sensors as ``IsaacContactSensor``, ``IsaacImuSensor``,
``IsaacJointStateSensor``, or ``IsaacRaycastSensor`` prims. These types derive from
``OmniSensor`` and include their matching model API. Each model API can only apply to its
corresponding sensor type. The shared ``IsaacPhysicsSensorAPI`` can apply to any of the
four physics sensor types and includes ``OmniSensorAPI``, which supplies the rational
``omni:sensor:frameRate``. A zero numerator requests a measurement on every evaluation.

The contact API supplies force thresholds, contact radius, and display color. The IMU API
supplies rolling-average filter widths. The joint state API supplies no properties: the
sensor reads the articulation that is the parent of its prim. The raycast API supplies
per-ray origins, directions, time offsets, range limits, and the output frame. Distances
use stage length units. Time offsets use seconds. Ray origins and directions use the
sensor's local coordinate frame.

The package does not define camera, RTX lidar, or RTX radar schemas. Deprecated
range, generic, and light-beam schemas are not provided.

Existing assets using ``IsaacContactSensor``, ``IsaacImuSensor``, or
``IsaacRaycastSensor`` remain recognized. These concrete types derive from
``OmniSensor`` and include the matching physics API, so inherited properties and
schema defaults resolve without adding API memberships to the asset. Batched
authoring creates these same concrete types.

Set the rational frame rate explicitly to preserve an asset's sampling frequency. The schemas do
not define the ``sensorPeriod`` attribute of earlier contact and IMU schemas or the ``enabled``
attribute of the earlier shared API. Assets that author them still load, but nothing reads them:
``omni:sensor:frameRate`` sets the sampling frequency, and ``isaac:sensor:enabled`` of the sensor's
RenderProduct decides whether a sensor participant serves it. The Isaac Sim 7.0 migration audit
flags them.

For batched authoring, use :ref:`isaacsim-client-prims-physics-sensors`. The standalone
schema package does not depend on those APIs.
The CMake package group is ``isaacsim_physics_sensor_schema``. Native resources
install under ``share/isaacsim/schemas/isaacsim_physics_sensor_schema``. Register
both the ``dependencies/omni_sensors`` and ``sensor_schema`` plugin directories
before using the schema registry in a native USD application.
