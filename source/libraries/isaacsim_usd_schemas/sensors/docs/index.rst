.. SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
.. SPDX-License-Identifier: Apache-2.0

.. _isaacsim-sensors-schema-library:

isaacsim-sensors-schema
=======================

The ``isaacsim-sensors-schema`` distribution provides shared capture and publication schemas.
Import its helpers from ``isaacsim.sensors.schema``. The CMake group is ``isaacsim_sensors_schema``.
It does not depend on sensor models, implementations, or the simulation participant.

Physics sensor configuration belongs to the separate ``isaacsim-physics-sensor-schema`` package,
imported as ``isaacsim.sensors.physics.schema``. Those schemas define IMU, contact, joint state, and raycast
configuration and use upstream OmniSensor properties for shared settings such as frame rate.
A scene can use both packages. RTX publication does not require the physics sensor schemas.

Publication configuration
-------------------------

``IsaacSensorPublicationAPI`` stores capture configuration on a prim.
The schema has three attributes:

.. list-table::
   :header-rows: 1

   * - Attribute
     - Type
     - Meaning
   * - ``isaac:sensor:enabled``
     - ``bool``
     - Enables capture when a consumer honors this setting. The default is ``true``.
   * - ``isaac:sensor:host``
     - ``uint``
     - Names the host whose sensor participant serves the sensor: a sensor participant serves the
       products whose host equals its own. The default is ``0``.
   * - ``isaac:sensor:provider``
     - ``token``
     - Names the token of the sensor participant provider that serves the sensor, such as a
       renderer's ``RENDERER_ID``. The schema defines no default value.

``isaacsim.sensors.schema`` names the schema and its attributes: ``SENSOR_SCHEMA``,
``ENABLED_ATTRIBUTE``, ``HOST_ATTRIBUTE`` and ``PROVIDER_ATTRIBUTE``.

The schema does not restrict prim types or start sensor capture.
Both Isaac Sim USD backends register the schema automatically.

To apply the schema to render products and author its attributes in batches, see
:ref:`isaacsim-client-prims-render-authoring`. The standalone schema package does not depend on
those APIs.

For standalone OpenUSD, register the resource path before importing ``pxr``:

.. literalinclude:: snippets/standalone_openusd.py
   :language: python
   :start-after: # [start-register]
   :end-before: # [end-register]
